package org.carlmontrobotics.lib199;

import java.io.Serializable;

import com.ctre.phoenix.ErrorCode;

import org.mockito.Mockito;
import org.mockito.invocation.InvocationOnMock;
import org.mockito.stubbing.Answer;

public class ErrorCodeAnswer implements Answer<Object>, Serializable {

    private static final long serialVersionUID = -4964720958493493935L;

    @Override
    public Object answer(InvocationOnMock invocation) throws Throwable {
        return invocation.getMethod().getReturnType() == ErrorCode.class
                ? ErrorCode.OK : Mockito.RETURNS_SMART_NULLS.answer(invocation);
    }
    
}
