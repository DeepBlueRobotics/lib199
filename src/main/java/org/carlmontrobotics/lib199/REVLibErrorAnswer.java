package org.carlmontrobotics.lib199;

import java.io.Serializable;

import com.revrobotics.REVLibError;

import org.mockito.Mockito;
import org.mockito.invocation.InvocationOnMock;
import org.mockito.stubbing.Answer;

public class REVLibErrorAnswer implements Answer<Object>, Serializable {

    private static final long serialVersionUID = -561160298532167923L;

    public static final REVLibErrorAnswer ANSWER = new REVLibErrorAnswer();

    @Override
    public Object answer(InvocationOnMock invocation) throws Throwable {
        return invocation.getMethod().getReturnType() == REVLibError.class
                ? REVLibError.kOk : Mockito.RETURNS_SMART_NULLS.answer(invocation);
    }
    
}
